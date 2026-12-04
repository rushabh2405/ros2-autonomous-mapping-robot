#!/usr/bin/env python3
"""ROS 2 Jazzy headless dashboard with mutually exclusive managed stacks."""
import argparse, base64, hmac, json, math, re, secrets, shutil, signal, struct, subprocess, threading, time, zlib, os
from pathlib import Path
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from array import array
from urllib.parse import urlsplit
from manager import Stack, NAV_NODES, ROBOT_NODES
import ssl, hashlib

ROOT = Path.home() / 'robot_ws'
MAPS = Path.home() / 'maps'
RADIUS, TRACK = .03409, .2391
NAME = re.compile(r'[A-Za-z0-9][A-Za-z0-9_-]{0,79}\Z')

def map_file(name):
    if not isinstance(name,str) or not NAME.fullmatch(name): raise ValueError('Invalid map name')
    p = MAPS / (name + '.yaml')
    if not p.is_file() or p.resolve().parent != MAPS.resolve(): raise ValueError('Map not found')
    return p

def png(w,h,rows):
    def chunk(t,d): return struct.pack('>I',len(d))+t+d+struct.pack('>I',zlib.crc32(t+d)&0xffffffff)
    return b'\x89PNG\r\n\x1a\n'+chunk(b'IHDR',struct.pack('>IIBBBBB',w,h,8,0,0,0,0))+chunk(b'IDAT',zlib.compress(b''.join(b'\0'+r for r in rows),3))+chunk(b'IEND',b'')

def grid_data(msg, version):
    w,h=msg.info.width,msg.info.height
    if not 0<w*h<=4_000_000: raise ValueError('Map size exceeds limit')
    lut=bytes([round(255*(1-min(i,100)/100)) for i in range(128)]+[128]*128)
    raw=bytes(array('b',msg.data)).translate(lut)
    o=msg.info.origin
    return dict(version=version,width=w,height=h,res=msg.info.resolution,origin=[o.position.x,o.position.y,yaw(o.orientation)],image='data:image/png;base64,'+base64.b64encode(png(w,h,(raw[j*w:(j+1)*w] for j in range(h-1,-1,-1)))).decode())

def yaw(q): return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))

def saved_preview(name):
    import yaml
    p=map_file(name); d=yaml.safe_load(p.read_text()); f=(p.parent/d['image']).resolve()
    if f.parent!=MAPS.resolve() or not f.is_file() or f.stat().st_size>12_000_000: raise ValueError('Unsupported map image')
    b=f.read_bytes()
    if f.suffix.lower() in ('.png','.jpg','.jpeg'):
        mime='png' if f.suffix.lower()=='.png' else 'jpeg'; data=b
    else:
        # Nav2 P5 PGM, including header comments. Do not strip binary pixels.
        m=re.match(rb'P5\s+(?:#[^\n]*\n\s*)*(\d+)\s+(?:#[^\n]*\n\s*)*(\d+)\s+(?:#[^\n]*\n\s*)*255(?:\r\n|\s)',b)
        if not m: raise ValueError('Expected 8-bit binary PGM or PNG/JPEG')
        w,h=map(int,m.groups()); raw=b[m.end():]
        if not 0<w*h<=4_000_000 or len(raw)!=w*h: raise ValueError('Invalid map image')
        data=png(w,h,(raw[j*w:(j+1)*w] for j in range(h))); mime='png'
    return dict(image='data:image/'+mime+';base64,'+base64.b64encode(data).decode(),res=d['resolution'],origin=d['origin'])

def delete_map(name):
    import yaml
    p=map_file(name); root=MAPS.resolve(); d=yaml.safe_load(p.read_text()); image=(root/d['image']).resolve()
    if image.parent!=root or image==p.resolve() or image.suffix.lower() not in ('.pgm','.png','.jpg','.jpeg'): raise ValueError('Unsafe map image reference')
    shared=False
    for other in MAPS.glob('*.yaml'):
        if other==p: continue
        try:
            data=yaml.safe_load(other.read_text()); shared|=(root/data['image']).resolve()==image
        except Exception: shared=True
    files=[p]+([] if shared else [image])+[root/(name+ext) for ext in ('.posegraph','.data')]
    # Remove YAML first so partial failures do not leave a selectable broken map.
    for f in files:
        if f.is_symlink(): raise ValueError('Refusing symlink deletion')
    for f in files: f.unlink(missing_ok=True)

def twist_for(x,y,rpm):
    limit=rpm*2*math.pi*RADIUS/60; v=y*limit; w=(-x if y>=0 else x)*min(1.05,2*limit/TRACK)
    peak=max(abs(v-w*TRACK/2),abs(v+w*TRACK/2)); scale=min(1,limit/peak) if peak else 1
    return v*scale,w*scale

class Manual:
    def __init__(self,cap): self.lock=threading.Lock(); self.cap=cap; self.ready=False; self.lease=None; self.deadline=0; self.seq=-1; self.v=self.w=0.; self.reason="Disarmed"
    def clear(self,reason="Disarmed"): self.lease=None; self.seq=-1; self.v=self.w=0.; self.reason=reason
    def expire(self):
        if self.lease and time.monotonic()>=self.deadline: self.clear("Motion heartbeat expired" if self.v or self.w else "Idle heartbeat expired")
    def arm(self):
        with self.lock:
            self.expire()
            if not self.ready or self.lease: raise ValueError('Manual mode not ready or already armed')
            self.lease=secrets.token_urlsafe(24); self.deadline=time.monotonic()+1.5; self.reason="Armed"; return self.lease
    def drive(self,d):
        x,y,rpm=(float(d[k]) for k in ('x','y','rpm')); seq=d['seq']
        if not all(map(math.isfinite,(x,y,rpm))) or not(-1<=x<=1 and -1<=y<=1 and 30<=rpm<=self.cap) or type(seq)!=int: raise ValueError('Invalid command')
        with self.lock:
            self.expire()
            if not self.ready or not self.lease or d.get('lease')!=self.lease or seq<=self.seq: raise ValueError(self.reason if not self.lease else "Stale command or wrong lease")
            self.seq=seq; self.v,self.w=twist_for(x,y,rpm); self.deadline=time.monotonic()+(.30 if self.v or self.w else 1.5)
    def stop(self):
        with self.lock: self.clear()

class Robot:
    def __init__(self,args):
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
        from geometry_msgs.msg import Twist, PoseWithCovarianceStamped
        from nav_msgs.msg import OccupancyGrid, Odometry, Path as RosPath
        from sensor_msgs.msg import LaserScan
        from nav2_msgs.action import NavigateToPose
        from nav2_msgs.srv import LoadMap
        from std_srvs.srv import Empty
        from lifecycle_msgs.srv import GetState
        from action_msgs.srv import CancelGoal
        from action_msgs.msg import GoalStatusArray
        from rcl_interfaces.srv import GetParameters
        from rclpy.action import ActionClient
        from tf2_ros import Buffer, TransformListener
        self.rclpy=rclpy; self.node=Node('robot_web_dashboard'); self.mode="idle"; self.manual=Manual(args.max_rpm); self.op=threading.RLock(); self.stack=Stack(ROOT); self.phase="Idle"; self.transition=False; self.nav_ready=False; self.life={}; self.last_life=0.; self.feedback=None; self.goal_started=0.; self.pub=None; self.life_pending={}; self.GetState=GetState
        self.Twist=Twist; self.Pose=PoseWithCovarianceStamped; self.Navigate=NavigateToPose; self.Load=LoadMap; self.Cancel=CancelGoal; self.GetParameters=GetParameters
        self.map=None; self.grid=None; self.version=0; self.odom=None; self.odom_at=0.; self.scan=None; self.scan_at=0.; self.points=[]; self.path=[]; self.path_at=0.; self.pose=None; self.amcl_at=0.; self.amcl_msg=None; self.init_at=0.; self.selected=None; self.goal_status='Idle'; self.goal_active=False; self.external_active=False; self.explorer=None; self.blocked=False; self.closed=False; self.shutting=False; self.map_snapshot=(None,0)
        n=self.node; q=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
        n.create_subscription(Odometry,'/odom',self.on_odom,10)
        n.create_subscription(OccupancyGrid,'/map',self.on_map,q); n.create_subscription(LaserScan,'/scan',self.on_scan,qos_profile_sensor_data)
        n.create_subscription(RosPath,'/plan',self.on_path,10)
        n.create_subscription(PoseWithCovarianceStamped,'/amcl_pose',self.on_amcl,q)
        n.create_subscription(GoalStatusArray,'/navigate_to_pose/_action/status',self.on_status,q)
        self.tf=Buffer(); self.listener=TransformListener(self.tf,n)
        self.nav=ActionClient(n,NavigateToPose,'/navigate_to_pose'); self.loader=n.create_client(LoadMap,'/map_server/load_map'); self.cancel=n.create_client(CancelGoal,'/navigate_to_pose/_action/cancel_goal'); self.params=n.create_client(GetParameters,'/amcl/get_parameters'); self.initial=n.create_publisher(PoseWithCovarianceStamped,'/initialpose',10)
        self.Empty=Empty; self.nomotion=n.create_client(Empty,'/request_nomotion_update')
        n.create_timer(.25,self.update_pose)
        self.life_clients={name:n.create_client(GetState,'/'+name+'/get_state') for name in (*NAV_NODES,'amcl','map_server')}
        n.create_timer(.05,self.manual_tick)
        n.create_timer(.5,self.lifecycle_tick)
    def lifecycle_tick(self):
        if self.mode not in ('navigation','mapping'): return
        required=(*NAV_NODES,'map_server','amcl') if self.mode=='navigation' else NAV_NODES
        for name in required:
            c=self.life_clients[name]; old=self.life_pending.get(name)
            if old and not old.done(): continue
            if not c.service_is_ready(): self.life[name]=('unavailable',0.); continue
            f=c.call_async(self.GetState.Request()); self.life_pending[name]=f
            def result(f,name=name):
                if self.life_pending.get(name) is not f: return
                try: self.life[name]=(f.result().current_state.label,time.monotonic())
                except Exception: self.life[name]=('error',0.)
            f.add_done_callback(result)
        self.nav_ready=self.lifecycle_ok(required) and self.stack.alive() and self.pose is not None and getattr(self,'tf_fresh',False) and time.monotonic()-self.scan_at<1.5 and time.monotonic()-self.odom_at<.6
    def lifecycle_ok(self,names):
        now=time.monotonic()
        return all(self.life.get(n,('',0))[0]=='active' and now-self.life.get(n,('',0))[1]<2.5 for n in names)
    def require_nav_ready(self):
        if not self.nav_ready or not self.lifecycle_ok((*NAV_NODES,'map_server','amcl') if self.mode=='navigation' else NAV_NODES): raise ValueError('Nav2 not ready: '+', '.join(n+': '+self.life.get(n,('waiting',0))[0] for n in NAV_NODES))
    def wait_until(self,fn,label,seconds=30):
        end=time.monotonic()+seconds
        while time.monotonic()<end and not self.shutting:
            if not self.stack.alive(): raise ValueError('Process exited: '+', '.join(self.stack.failures())+'; see web_control/logs')
            if fn(): return
            time.sleep(.15)
        raise ValueError('Timed out waiting for '+label+'; see web_control/logs')
    def reset_data(self):
        self.map=self.grid=None; self.map_snapshot=(None,self.version); self.pose=None; self.scan=None; self.odom=None; self.odom_at=self.scan_at=self.amcl_at=self.init_at=0.; self.selected=None; self.path=[]; self.points=[]; self.amcl_msg=None; self.goal_active=self.external_active=False; self.blocked=False; self.nav_ready=False; self.life.clear(); self.goal_status='Idle'; self.feedback=None; self.goal_started=0.
        for f in self.life_pending.values(): f.cancel()
        self.life_pending.clear(); self.tf.clear()
    def stop_stack(self):
        self.manual.stop()
        if self.mode in ('mapping','navigation'):
            try: self.stop()
            except Exception as e: print('Cancellation before shutdown:',e,flush=True)
        with self.manual.lock:
            pub=self.pub; self.pub=None; self.manual.ready=False
            if pub is not None: pub.publish(self.Twist())
        if pub is not None: time.sleep(.2); self.node.destroy_publisher(pub)
        self.stack.stop(); self.mode='idle'; self.reset_data()
        if not self.shutting: self.wait_until(lambda:not (self.names() & (ROBOT_NODES-{'robot_web_dashboard'})),'old ROS nodes to exit',15)
        self.manual.ready=False
    def switch(self,mode,name=None):
        if mode not in ('idle','manual','mapping','navigation'): raise ValueError('Invalid mode')
        path=map_file(name) if mode=='navigation' else None
        if path: saved_preview(name)
        if self.transition or self.shutting: raise ValueError('Mode transition unavailable')
        if mode!='idle' and (self.goal_active or self.external_active or (self.explorer and self.explorer.poll() is None)): raise ValueError('Stop active navigation or exploration first')
        self.transition=True
        try:
            self.phase='Stopping old mode'; self.stop_stack()
            if mode=='idle': self.phase='Idle'; return
            self.phase='Starting '+mode; self.mode=mode; self.stack.base(mode)
            self.wait_until(lambda:'motor_bridge' in self.names() and time.monotonic()-self.odom_at<.6,'motor bridge and odometry')
            if mode=='manual':
                self.pub=self.node.create_publisher(self.Twist,'/cmd_vel',10); self.phase='Manual ready; arm to drive'; return
            self.wait_until(lambda:time.monotonic()-self.scan_at<1.5,'LiDAR')
            if mode=='navigation':
                self.stack.localization(path)
                self.wait_until(lambda:self.lifecycle_ok(('map_server','amcl')) and self.grid is not None,'map server and AMCL')
                self.selected=name; self.phase='Set initial pose; Nav2 starts after localization'; return
            self.stack.slam(); self.wait_until(lambda:self.grid is not None and self.pose is not None and getattr(self,'tf_fresh',False),'SLAM map and transform',45)
            self.stack.nav(mode); self.phase='Waiting for Nav2'; self.wait_until(lambda:self.nav_ready,'Nav2 activation',60); self.phase='Exploration ready'
        except Exception as e:
            try: self.stop_stack()
            except Exception as stop_error: self.blocked=True; self.phase='STOP FAILED: '+str(stop_error); raise
            self.phase='Startup failed: '+str(e); raise
        finally: self.transition=False
    def start_navigation_after_pose(self):
        self.transition=True
        try: self._start_navigation_after_pose()
        except Exception as e: self.phase='Nav2 startup failed: '+str(e); raise
        finally: self.transition=False
    def _start_navigation_after_pose(self):
        self.phase='Waiting for fresh AMCL pose and transform'
        if not self.init_at: raise ValueError('Set initial pose first')
        next_request=0.; pending=None
        def localized():
            nonlocal next_request,pending
            now=time.monotonic()
            checks={'new AMCL pose':self.amcl_at>self.init_at,'map transform':self.pose is not None and getattr(self,'tf_fresh',False),'LiDAR':now-self.scan_at<1.5,'odometry':now-self.odom_at<.6,'AMCL/map server active':self.lifecycle_ok(('amcl','map_server'))}
            missing=[k for k,v in checks.items() if not v]
            self.phase='Waiting for: '+', '.join(missing) if missing else 'Localization ready'
            if not missing: return True
            if now>=next_request and (pending is None or pending.done()):
                next_request=now+1.0
                if self.nomotion.service_is_ready():
                    pending=self.nomotion.call_async(self.Empty.Request())
            return False
        try:
            self.wait_until(localized,'initial localization',30)
        except ValueError as e:
            raise ValueError(str(e)+'; '+self.phase) from e
        if 'nav2' in self.stack.jobs and not self.nav_ready:
            self.stack.stop_names(['nav2']); self.life={k:v for k,v in self.life.copy().items() if k not in NAV_NODES}; self.nav_ready=False
            self.wait_until(lambda:not (self.names() & set(NAV_NODES)),'old Nav2 nodes to exit',15)
        if 'nav2' not in self.stack.jobs: self.stack.nav('navigation')
        self.phase='Waiting for Nav2 activation'; self.wait_until(lambda:self.nav_ready,'Nav2 activation',60); self.phase='Navigation ready'
    def names(self): return {name for name,ns in self.node.get_node_names_and_namespaces()}
    def on_odom(self,m): self.odom=m; self.odom_at=time.monotonic()
    def on_scan(self,m): self.scan=m; self.scan_at=time.monotonic()
    def on_path(self,m): self.path=[[p.pose.position.x,p.pose.position.y] for p in m.poses[::max(1,len(m.poses)//400)]] if m.header.frame_id=='map' else []; self.path_at=time.monotonic()
    def on_amcl(self,m):
        self.amcl_msg=m
        if self.init_at and (m.header.stamp.sec*1000000000+m.header.stamp.nanosec)<getattr(self,'init_stamp',0): return
        self.amcl_at=time.monotonic()
    def on_status(self,m): self.external_active=any(s.status in (1,2,3) for s in m.status_list)
    def on_map(self,m):
        if self.mode not in ('mapping','navigation'): return
        self.grid=m; self.version+=1; self.map_snapshot=(m,self.version); self.map=None
    def update_pose(self):
        from rclpy.time import Time
        try:
            t=self.tf.lookup_transform('map','base_link',Time()); self.pose=[t.transform.translation.x,t.transform.translation.y,yaw(t.transform.rotation)]; age=(self.node.get_clock().now().nanoseconds-(t.header.stamp.sec*1000000000+t.header.stamp.nanosec))/1e9; self.tf_fresh=abs(age)<2.0
        except Exception: self.pose=None; self.tf_fresh=False
        self.points=[]
        if self.scan is not None and time.monotonic()-self.scan_at<1.5:
            try:
                scan=self.scan; t=self.tf.lookup_transform('map',scan.header.frame_id,Time()); x,y,a=t.transform.translation.x,t.transform.translation.y,yaw(t.transform.rotation)
                for i in range(0,len(scan.ranges),max(1,len(scan.ranges)//180)):
                    r=scan.ranges[i]; angle=a+scan.angle_min+i*scan.angle_increment
                    if math.isfinite(r) and scan.range_min<=r<=min(scan.range_max,8.): self.points.append([x+r*math.cos(angle),y+r*math.sin(angle)])
            except Exception: self.points=[]
    def manual_tick(self):
        if self.mode!="manual" or self.pub is None: return
        n=self.node; conflict=n.count_publishers('/cmd_vel')>1 or bool(self.names() & {'controller_server','collision_monitor','house_explorer','bt_navigator'})
        with self.manual.lock:
            if self.pub is None or self.mode!='manual': return
            self.manual.ready=not self.shutting and not self.transition and self.stack.alive() and not conflict and 'motor_bridge' in self.names() and time.monotonic()-self.odom_at<.6 and n.count_subscribers('/cmd_vel')>0
            if not self.manual.ready and self.manual.lease: self.manual.clear("ROS conflict or stale odometry")
            self.manual.expire(); msg=self.Twist(); msg.linear.x=self.manual.v; msg.angular.z=self.manual.w
            if not conflict: self.pub.publish(msg)
    def wait(self,f,seconds=6):
        done=threading.Event(); f.add_done_callback(lambda _:done.set())
        if not done.wait(seconds): raise ValueError('ROS request timed out; use physical cutoff if movement continues')
        return f.result()
    def service(self,client,req,seconds=6):
        if not client.wait_for_service(timeout_sec=.5): raise ValueError('Required ROS service unavailable')
        return self.wait(client.call_async(req),seconds)
    def require(self,mode):
        if self.closed or self.shutting or self.transition or self.mode!=mode: raise ValueError('Start dashboard in '+mode+' mode')
    def idle(self):
        if self.blocked or self.goal_active or self.external_active or 'house_explorer' in self.names() or (self.explorer and self.explorer.poll() is None): raise ValueError('Stop active goals/exploration first; restart if cancel failed')
        if time.monotonic()-self.odom_at>.6: raise ValueError('No fresh odometry')
        t=self.odom.twist.twist
        if abs(t.linear.x)>.03 or abs(t.angular.z)>.1: raise ValueError('Robot must be stationary')
    def valid_point(self,d):
        if d.get('name')!=self.selected or d.get('version')!=self.version: raise ValueError('Map changed; select a fresh point')
        x,y,a=(float(d[k]) for k in ('x','y','yaw'))
        if not all(map(math.isfinite,(x,y,a))) or abs(a)>math.pi+1e-6 or self.grid is None: raise ValueError('Invalid pose or no map')
        m=self.grid; o=m.info.origin; th=yaw(o.orientation); dx=x-o.position.x; dy=y-o.position.y; c,s=math.cos(th),math.sin(th)
        i=math.floor((c*dx+s*dy)/m.info.resolution); j=math.floor((-s*dx+c*dy)/m.info.resolution)
        if not(0<=i<m.info.width and 0<=j<m.info.height) or not 0<=m.data[j*m.info.width+i]<50: raise ValueError('Select a free cell in the live map')
        return x,y,a
    def fill(self,p,xyz):
        x,y,a=xyz; p.position.x=x; p.position.y=y; p.orientation.z=math.sin(a/2); p.orientation.w=math.cos(a/2)
    def stop(self):
        if self.mode in ('idle','manual'): self.manual.stop(); return
        # Stop the owned explorer first, then cancel all NavigateToPose goals.
        if self.explorer and self.explorer.poll() is None:
            os.killpg(self.explorer.pid,signal.SIGINT)
            try: self.explorer.wait(timeout=3)
            except subprocess.TimeoutExpired:
                os.killpg(self.explorer.pid,signal.SIGTERM)
                try: self.explorer.wait(timeout=2)
                except subprocess.TimeoutExpired: os.killpg(self.explorer.pid,signal.SIGKILL); self.explorer.wait(timeout=2)
        self.explorer=None
        if 'house_explorer' in self.names():
            # An external explorer cannot be stopped safely by this dashboard.
            self.blocked=True
            if self.cancel.service_is_ready(): self.service(self.cancel,self.Cancel.Request())
            raise ValueError('Explorer still present; stop its original terminal and use physical cutoff if needed')
        if self.cancel.service_is_ready():
            try:
                res=self.service(self.cancel,self.Cancel.Request())
                if res.return_code not in (0,3): raise ValueError('Cancel rejected')
                self.goal_status='Cancel requested; verify robot stopped'
            except Exception: self.blocked=True; raise
        elif self.goal_active or self.external_active: self.blocked=True; raise ValueError('Cannot cancel; use physical motor cutoff')
    def command(self,route,d):
        if route=='disarm':
            with self.manual.lock:
                if d.get('lease') and d['lease']==self.manual.lease: self.manual.clear('Operator disarmed')
            return {}
        if route=='drive': self.require('manual'); self.manual.drive(d); return {}
        if route=='arm':
            if not _DIAG_LOCK.acquire(blocking=False): raise ValueError('Wait for the diagnostic command to finish')
            try: self.require('manual'); return {'lease':self.manual.arm()}
            finally: _DIAG_LOCK.release()
        if route=='stop' and self.mode=='manual': self.manual.stop(); return {}
        with self.op:
            if route=='switch':
                self.switch(d.get('mode'),d.get('name')); return {'message':self.phase}
            if route=='delete':
                if self.transition or self.mode=='navigation': raise ValueError('Stop navigation mode before deleting maps')
                if d.get('confirmed') is not True: raise ValueError('Confirm map deletion')
                delete_map(d.get('name')); return {'message':'Map deleted'}
            if route=='retry':
                self.require('navigation'); self.idle(); self.start_navigation_after_pose(); return {'message':self.phase}
            if route=='stop': self.stop(); return {}
            if self.closed or self.shutting: raise ValueError('Server shutting down')
            if route=='load':
                self.require('navigation'); self.idle(); p=map_file(d['name']); saved_preview(d['name'])
                req=self.GetParameters.Request(); req.names=['first_map_only']; r=self.service(self.params,req)
                if not r.values or r.values[0].type!=1 or r.values[0].bool_value: raise ValueError('AMCL must accept new maps (first_map_only=false)')
                self.selected=None; self.init_at=0.; self.path=[]; self.amcl_at=0.; req=self.Load.Request(); req.map_url=str(p); old=self.version
                res=self.service(self.loader,req,15)
                if res.result!=0: raise ValueError('Map server rejected map')
                end=time.monotonic()+4
                while self.version<=old and time.monotonic()<end: time.sleep(.05)
                if self.version<=old: raise ValueError('No new /map received')
                self.selected=d['name']; self.goal_status='Map loaded. Set initial pose.'; return {}
            if route=='pose':
                self.require('navigation'); self.idle()
                if not self.selected or self.node.count_subscribers('/initialpose')<1: raise ValueError('Load map and wait for AMCL first')
                m=self.Pose(); m.header.frame_id='map'; m.header.stamp=self.node.get_clock().now().to_msg(); self.fill(m.pose.pose,self.valid_point(d)); m.pose.covariance[0]=.25; m.pose.covariance[7]=.25; m.pose.covariance[35]=.0685; self.init_stamp=m.header.stamp.sec*1000000000+m.header.stamp.nanosec; self.init_at=time.monotonic(); self.amcl_at=0.; self.initial.publish(m); self.start_navigation_after_pose(); return {'message':self.phase}
            if route=='goal':
                self.require('navigation'); self.idle()
                if not self.selected or not self.init_at or self.amcl_at<=self.init_at or self.pose is None or time.monotonic()-self.scan_at>1.5: raise ValueError('Load map, set initial pose and wait for AMCL/LiDAR')
                if d.get('confirmed') is not True: raise ValueError('Confirm localization and clear operating area')
                self.require_nav_ready()
                if not self.nav.wait_for_server(timeout_sec=.5): raise ValueError('Nav2 unavailable')
                g=self.Navigate.Goal(); g.pose.header.frame_id='map'; g.pose.header.stamp=self.node.get_clock().now().to_msg(); self.fill(g.pose.pose,self.valid_point(d)); self.goal_active=True; self.goal_status='Sending goal'; self.goal_started=time.monotonic(); self.feedback=None
                try: handle=self.wait(self.nav.send_goal_async(g,feedback_callback=lambda f:setattr(self,"feedback",f.feedback)))
                except Exception: self.blocked=True; raise
                if not handle.accepted: self.goal_active=False; self.goal_status='Rejected'; raise ValueError('Nav2 rejected goal')
                self.goal_status='Navigating'; handle.get_result_async().add_done_callback(self.finished); return {}
            if route=='explore':
                self.require('mapping'); self.idle()
                if self.grid is None or self.pose is None or time.monotonic()-self.scan_at>1.5 or not self.nav.server_is_ready() or 'collision_monitor' not in self.names(): raise ValueError('Wait for SLAM, LiDAR and Nav2')
                self.require_nav_ready()
                self.explorer=subprocess.Popen(['ros2','run','motor_bridge','explorer','--ros-args','-p','enable_navigation:=true'],cwd=ROOT,start_new_session=True); return {}
            if route=='save':
                self.require('mapping'); self.idle(); name=d.get('name')
                if self.grid is None or not isinstance(name,str) or not NAME.fullmatch(name): raise ValueError('Enter a valid map name')
                MAPS.mkdir(exist_ok=True); p=MAPS/name
                if any(MAPS.glob(name+'.*')): raise ValueError('Map already exists')
                r=subprocess.run(['ros2','run','nav2_map_server','map_saver_cli','-f',str(p),'--ros-args','-p','save_map_timeout:=10.0'],timeout=25,capture_output=True,text=True)
                if r.returncode or not p.with_suffix('.yaml').exists(): raise ValueError('Map save failed: '+r.stderr[-300:])
                try:
                    result=subprocess.run(['ros2','service','call','/slam_toolbox/serialize_map','slam_toolbox/srv/SerializePoseGraph',json.dumps({'filename':str(p)})],timeout=15,capture_output=True,text=True)
                    serialized=result.returncode==0 and p.with_suffix('.posegraph').is_file() and p.with_suffix('.data').is_file()
                except subprocess.TimeoutExpired: serialized=False
                return {'message':'Map and SLAM session saved.' if serialized else 'YAML/image saved. SLAM posegraph not confirmed; navigation map is usable.'}
            raise ValueError('Unknown operation')
    def finished(self,f):
        try: self.goal_status={4:'Goal reached',5:'Cancelled',6:'Goal failed'}.get(f.result().status,'Finished')
        except Exception: self.goal_status='Action error'
        self.goal_active=False
    # BEGIN COMPACT OVERVIEW
    def overview_status(self):
        # Read-only monitoring, cached separately from motor control. No ROS CLI or subprocesses.
        now = time.monotonic()
        mode = self.mode
        cached = getattr(self, '_overview_cache', None)
        if cached and cached[0] == mode and now - cached[1] < 2.0:
            return cached[2]
        result = {'ram_used': None, 'ram_total': None, 'uptime': None, 'components': {}}
        try:
            mem = {line.split(':', 1)[0]: int(line.split()[1]) for line in Path('/proc/meminfo').read_text().splitlines() if line.startswith(('MemTotal:', 'MemAvailable:'))}
            result['ram_total'] = round(mem['MemTotal'] / 1048576, 2)
            result['ram_used'] = round((mem['MemTotal'] - mem['MemAvailable']) / 1048576, 2)
        except (OSError, ValueError, KeyError, IndexError): pass
        try: result['uptime'] = float(Path('/proc/uptime').read_text().split()[0])
        except (OSError, ValueError, IndexError): pass
        c = result['components']
        def put(key, label, tone): c[key] = {'label': label, 'tone': tone}
        def waiting(key, label='Waiting'):
            put(key, 'Starting' if self.transition else label, 'warn')
        def standby(key, present=False):
            put(key, 'Unexpected node' if present else 'Standby', 'warn' if present else 'off')
        put('pi', 'Online', 'ok')
        try: names = self.names()
        except Exception:
            for key in ('motor','lidar','tf','slam','mapserver','amcl','nav2'): put(key,'Unknown','off')
            return result
        moving_mode = mode in ('manual','mapping','navigation')
        auto = mode in ('mapping','navigation')
        motor = 'motor_bridge' in names
        odom = self.odom is not None and now - self.odom_at < .6
        if not moving_mode: standby('motor', motor)
        elif motor and odom: put('motor','Feedback received','ok')
        else: waiting('motor','No feedback' if motor else 'Unavailable')
        lidar = bool(names & {'sllidar_node','rplidar_node','rplidar_composition'})
        scan = self.scan is not None and now - self.scan_at < 1.5
        if not auto: standby('lidar', lidar)
        elif scan: put('lidar','Active','ok')
        else: waiting('lidar','No scans')
        odom_tf = False
        if moving_mode and odom:
            try:
                from rclpy.time import Time
                t = self.tf.lookup_transform('odom','base_link',Time())
                stamp = t.header.stamp.sec * 1000000000 + t.header.stamp.nanosec
                age = (self.node.get_clock().now().nanoseconds - stamp) / 1e9
                odom_tf = abs(age) < 2.0
            except Exception: pass
        map_tf = self.pose is not None and getattr(self,'tf_fresh',False)
        if not moving_mode: standby('tf', motor)
        elif odom and odom_tf:
            if auto and not map_tf: waiting('tf','Waiting for map TF')
            else: put('tf','Active','ok')
        else: waiting('tf','No fresh odom / TF')
        slam = 'slam_toolbox' in names
        explorer = 'house_explorer' in names
        if mode != 'mapping': standby('slam', slam or explorer)
        elif slam and self.grid is not None and map_tf:
            put('slam','Exploring' if explorer and self.explorer and self.explorer.poll() is None else 'Mapping ready','ok')
        else: waiting('slam','Waiting for map' if slam else 'Unavailable')
        if mode != 'navigation':
            standby('mapserver','map_server' in names)
            standby('amcl','amcl' in names)
        else:
            if self.lifecycle_ok(('map_server',)) and self.grid is not None: put('mapserver','Active','ok')
            else: waiting('mapserver','Not ready')
            if self.lifecycle_ok(('amcl',)) and self.init_at and self.amcl_at > self.init_at and map_tf: put('amcl','Localized','ok')
            elif self.lifecycle_ok(('amcl',)): waiting('amcl','Awaiting initial pose / TF')
            else: waiting('amcl','Not ready')
        if not auto: standby('nav2',bool(names & set(NAV_NODES)))
        elif self.blocked: put('nav2','Blocked','fault')
        elif self.nav_ready and self.lifecycle_ok((*NAV_NODES,'map_server','amcl') if mode=='navigation' else NAV_NODES) and self.stack.alive() and odom and scan and map_tf:
            put('nav2','Ready','ok')
        else: waiting('nav2','Not ready')
        self._overview_cache = (mode, now, result)
        return result
    # END COMPACT OVERVIEW
    def status(self):
        now=time.monotonic(); odom=self.odom if now-self.odom_at<1.0 else None; v=w=None
        if odom: v=odom.twist.twist.linear.x; w=odom.twist.twist.angular.z
        try: temp=float(Path('/sys/class/thermal/thermal_zone0/temp').read_text())/1000
        except OSError: temp=None
        return dict(overview=self.overview_status(),phase=('Process exited: '+', '.join(self.stack.failures())+'; stop mode and inspect logs' if self.stack.failures() else self.phase),transition=self.transition,nav_ready=self.nav_ready,lifecycle={k:v[0] for k,v in self.life.copy().items()},manual_reason=self.manual.reason,speed=v,elapsed=(now-self.goal_started if self.goal_active and self.goal_started else None),remaining=(float(self.feedback.distance_remaining) if self.goal_active and self.feedback is not None and math.isfinite(self.feedback.distance_remaining) else None),mode=self.mode,ready=self.manual.ready,armed=bool(self.manual.lease),max_rpm=self.manual.cap,odom=odom is not None,rpm=None if v is None else v*60/(2*math.pi*RADIUS),left=None if v is None else (v-w*TRACK/2)*60/(2*math.pi*RADIUS),right=None if v is None else (v+w*TRACK/2)*60/(2*math.pi*RADIUS),temp=temp,free=shutil.disk_usage('/').free/2**30,scan=now-self.scan_at<1.5,pose=self.pose,points=self.points,path=self.path if now-self.path_at<3 else [],map_version=self.version,selected=self.selected,localized=bool(self.init_at and self.amcl_at>self.init_at and self.pose is not None),goal=self.goal_status,active=self.goal_active or self.external_active,exploring=bool(self.explorer and self.explorer.poll() is None),blocked=self.blocked)
    def live_map(self):
        msg,version=self.map_snapshot
        if msg is None: raise ValueError('Waiting for /map')
        if self.map is None or self.map['version']!=version: self.map=grid_data(msg,version)
        return self.map


# BEGIN DASHBOARD DIAGNOSTICS
_DIAG_LOCK = threading.Lock()
_DIAG_LAST = 0.0
_DIAG_COMMANDS = {
    'free -h': ['free', '-h'],
    'df -h /': ['df', '-h', '/'],
    'uptime': ['uptime'],
    'hostname -I': ['hostname', '-I'],
    'temperature': ['cat', '/sys/class/thermal/thermal_zone0/temp'],
    'ros2 node list': ['ros2', 'node', 'list', '--no-daemon'],
    'ros2 topic list': ['ros2', 'topic', 'list', '--no-daemon'],
    'ros2 action list': ['ros2', 'action', 'list'],
    'systemctl status robot-web': ['systemctl', 'status', 'robot-web', '--no-pager', '-l'],
    'journalctl -u robot-web': ['journalctl', '-u', 'robot-web', '-n', '60', '--no-pager', '-o', 'short-iso'],
    'ros2 lifecycle get /amcl': ['ros2', 'lifecycle', 'get', '/amcl'],
    'ros2 lifecycle get /bt_navigator': ['ros2', 'lifecycle', 'get', '/bt_navigator'],
    'ros2 lifecycle get /planner_server': ['ros2', 'lifecycle', 'get', '/planner_server'],
    'ros2 lifecycle get /controller_server': ['ros2', 'lifecycle', 'get', '/controller_server'],
    'ros2 lifecycle get /collision_monitor': ['ros2', 'lifecycle', 'get', '/collision_monitor'],
}
for _log in ('motor', 'lidar', 'description', 'amcl', 'map_server', 'localization', 'nav2', 'slam'):
    _DIAG_COMMANDS['log '+_log] = ['tail', '-c', '24000', str(ROOT/'web_control'/'logs'/(_log+'.log'))]

def diagnostic(robot, request):
    global _DIAG_LAST
    command = request.get('command')
    if not isinstance(command, str) or command not in _DIAG_COMMANDS:
        raise ValueError('Command not allowed. Use help to see the read-only commands.')
    if not _DIAG_LOCK.acquire(blocking=False):
        raise ValueError('A diagnostic command is already running.')
    # Share the operation lock with mode transitions, not the motor heartbeat.
    locked = False
    try:
        locked = robot.op.acquire(blocking=False)
        if not locked or robot.transition:
            raise ValueError('Wait for the current mode transition to finish.')
        if robot.manual.lease or robot.goal_active or robot.external_active or (robot.explorer and robot.explorer.poll() is None):
            raise ValueError('Stop driving, navigation or exploration before running diagnostics.')
        now = time.monotonic()
        if now - _DIAG_LAST < 1.0:
            raise ValueError('Wait one second before the next diagnostic command.')
        _DIAG_LAST = now
        env = dict(os.environ, SYSTEMD_PAGER='cat', SYSTEMD_COLORS='0', LC_ALL='C')
        try:
            result = subprocess.run(_DIAG_COMMANDS[command], cwd=ROOT, env=env,
                                    stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                                    stderr=subprocess.STDOUT, timeout=10, check=False)
            output = result.stdout.decode('utf-8', errors='replace')
            if command == 'temperature' and result.returncode == 0:
                try: output = f'{float(output.strip())/1000:.1f} C\n'
                except ValueError: pass
            return {'output': output[-24000:], 'exit_code': result.returncode}
        except subprocess.TimeoutExpired as e:
            output = (e.stdout or b'').decode('utf-8', errors='replace')[-23000:]
            return {'output': output + '\nDiagnostic timed out after 10 seconds.', 'exit_code': 124}
        except OSError as e:
            return {'output': str(e), 'exit_code': 1}
    finally:
        if locked: robot.op.release()
        _DIAG_LOCK.release()
# END DASHBOARD DIAGNOSTICS

def handler(robot,code):
    html=Path(__file__).with_name('index.html').read_bytes()
    class H(BaseHTTPRequestHandler):
        protocol_version='HTTP/1.1'
        def setup(self):
            self.request.settimeout(4)
            if getattr(self.server,'tls_context',None): self.request=self.server.tls_context.wrap_socket(self.request,server_side=True)
            super().setup()
        def log_message(self,*args): pass
        def reply(self,status,data,mime='application/json'):
            body=data if isinstance(data,bytes) else json.dumps(data,allow_nan=False).encode(); self.send_response(status); self.send_header('Content-Type',mime); self.send_header('Content-Length',str(len(body))); self.send_header('Cache-Control','no-store'); self.send_header('X-Content-Type-Options','nosniff'); self.send_header('X-Frame-Options','DENY'); self.send_header('Referrer-Policy','no-referrer'); self.end_headers()
            try: self.wfile.write(body)
            except OSError: pass
        def do_GET(self):
            if urlsplit(self.path).path in ('/','/index.html'): self.reply(200,html,'text/html; charset=utf-8')
            else: self.reply(404,{'error':'Not found'})
        def do_POST(self):
            if not hmac.compare_digest(hashlib.sha256(self.headers.get('X-Robot-Code','').encode()).digest(),code): time.sleep(.35); self.close_connection=True; self.reply(403,{'error':'Incorrect password'}); return
            try:
                n=int(self.headers.get('Content-Length','0'))
                if not 0<n<=4096: raise ValueError('Invalid request size')
                d=json.loads(self.rfile.read(n)); route=urlsplit(self.path).path.removeprefix('/api/')
                if not isinstance(d,dict): raise ValueError('Invalid request')
                if route=='status': out=robot.status()
                elif route=='maps': out={'maps':sorted(p.stem for p in MAPS.glob('*.yaml') if NAME.fullmatch(p.stem) and p.resolve().parent==MAPS.resolve())}
                elif route=='preview': out=saved_preview(d['name'])
                elif route=='map': out=robot.live_map()
                elif route=='diagnostic': out=diagnostic(robot,d)
                elif route in ('drive','arm','disarm') or (route=='stop' and robot.mode=='manual'): out=robot.command(route,d)
                else:
                    if not robot.op.acquire(blocking=False): raise ValueError('Another operation is in progress. Wait for readiness; use physical cutoff if necessary.')
                    try: out=robot.command(route,d)
                    finally: robot.op.release()
                self.reply(200,out)
            except Exception as e: self.reply(409,{'error':str(e)[:500]})
    return H

def main():
    p=argparse.ArgumentParser(); p.add_argument('--mode',default='idle',choices=['idle']); p.add_argument('--password-file',default=str(ROOT/'web_control/password.sha256')); p.add_argument('--tls-cert'); p.add_argument('--tls-key'); p.add_argument('--bind',default='127.0.0.1'); p.add_argument('--port',type=int,default=8080); p.add_argument('--max-rpm',type=int,choices=range(50,201),default=200); a=p.parse_args()
    import rclpy
    code=bytes.fromhex(Path(a.password_file).read_text().strip())
    if len(code)!=32: raise ValueError('Invalid password digest')
    if a.bind!='127.0.0.1' and not (a.tls_cert and a.tls_key): raise ValueError('TLS required for LAN access')
    rclpy.init(); robot=Robot(a); server=ThreadingHTTPServer((a.bind,a.port),handler(robot,code)); server.daemon_threads=True
    if a.tls_cert and a.tls_key:
        ctx=ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER); ctx.load_cert_chain(a.tls_cert,a.tls_key); server.tls_context=ctx
    worker=threading.Thread(target=server.serve_forever,daemon=True); worker.start()
    # Keep executor alive during shutdown cancellation. SIGTERM uses same path.
    quit_event=threading.Event(); signal.signal(signal.SIGINT,lambda *_:quit_event.set()); signal.signal(signal.SIGTERM,lambda *_:quit_event.set())
    def spin():
        while rclpy.ok() and not robot.closed: rclpy.spin_once(robot.node,timeout_sec=.1)
    executor=threading.Thread(target=spin,daemon=True); executor.start()
    print(f'Idle dashboard listening on {a.bind}:{a.port}',flush=True)
    if a.bind!='127.0.0.1': print('Use trusted private LAN only. Verify TLS certificate.',flush=True)
    try:
        while not quit_event.wait(.2) and rclpy.ok(): pass
    finally:
        robot.shutting=True; robot.manual.stop(); server.shutdown(); server.server_close()
        try:
            with robot.op: robot.stop_stack()
            time.sleep(.2)
        except Exception as e: print('Stop failed: use physical cutoff:',e,flush=True)
        robot.closed=True; executor.join(timeout=2); robot.node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
if __name__=='__main__': main()
