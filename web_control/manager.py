"""Own only the process groups started by this dashboard; no global pkill."""
import os, signal, subprocess, time
from pathlib import Path

NAV_NODES=('controller_server','planner_server','behavior_server','collision_monitor','bt_navigator')
ROBOT_NODES=set(NAV_NODES)|{'motor_bridge','amcl','map_server','slam_toolbox','house_explorer','robot_state_publisher','sllidar_node','rplidar_node','lifecycle_manager_navigation','lifecycle_manager_localization','robot_web_dashboard','twist_mux'}

class Stack:
    def __init__(self,root):
        self.root=root; self.jobs={}; self.logdir=root/'web_control'/'logs'; self.logdir.mkdir(parents=True,exist_ok=True)
    def start(self,name,*args):
        if name in self.jobs: raise ValueError(name+' already started')
        # bounded history: one truncated log per component per start
        with (self.logdir/(name+'.log')).open('w') as log:
            p=subprocess.Popen(args,cwd=self.root,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        self.jobs[name]=p
    def alive(self):
        return all(p.poll() is None for p in self.jobs.copy().values())
    def failures(self):
        return [name for name,p in self.jobs.copy().items() if p.poll() is not None]
    def nav_startup_error(self):
        # Read only this launch's bounded log tail; start() truncates old logs.
        if 'nav2' not in self.jobs: return None
        try:
            with (self.logdir/'nav2.log').open('rb') as log:
                log.seek(max(0, os.fstat(log.fileno()).st_size-65536))
                lines=log.read(65536).decode(errors='replace').splitlines()
        except OSError: return None
        for i,line in enumerate(lines):
            if 'Aborting bringup' in line or 'Failed to bring up all requested nodes' in line:
                detail=next((x.split(']: ',1)[-1] for x in reversed(lines[max(0,i-12):i]) if 'Failed to change state' in x), line.split(']: ',1)[-1])
                return 'Nav2 initialization failed: '+detail
        return None
    def stop_names(self,names):
        items=[(n,self.jobs[n]) for n in names if n in self.jobs]
        def group_alive(p):
            try: os.killpg(p.pid,0); return True
            except ProcessLookupError: return False
        for sig,delay in ((signal.SIGINT,3),(signal.SIGTERM,2),(signal.SIGKILL,1)):
            for _,p in items:
                if group_alive(p):
                    try: os.killpg(p.pid,sig)
                    except ProcessLookupError: pass
            end=time.monotonic()+delay
            while time.monotonic()<end:
                for _,p in items: p.poll()
                if not any(group_alive(p) for _,p in items): break
                time.sleep(.1)
        for n,p in items:
            p.poll()
            if group_alive(p): raise ValueError('Process group still present: '+n+'; use motor cutoff')
            self.jobs.pop(n,None)
    def stop(self): self.stop_names(list(self.jobs)[::-1])
    def base(self,mode):
        args=['ros2','run','motor_bridge','motor_bridge']
        if mode!='mapping': args+=['--ros-args','-p','min_rpm:=25.0','-p','allow_min_rpm_boost:=false']
        self.start('motor',*args)
        if mode!='manual':
            self.start('description','ros2','launch','robot_description','display.launch.py')
    def nav(self,mode):
        cfg=self.root/'config'/('nav2_params.yaml' if mode=='mapping' else 'nav2_navigation.yaml')
        if not cfg.is_file(): raise ValueError('Missing '+str(cfg))
        args=[]
        if mode=='mapping':
            self.start('mux','ros2','run','twist_mux','twist_mux','--ros-args','--params-file',str(self.root/'config/mapping_mux.yaml'),'-r','cmd_vel_out:=/cmd_vel_nav')
            args=['auto_velocity_topic:=cmd_vel_auto']
        self.start('nav2','ros2','launch',str(self.root/'launch/navigation_no_docking.launch.py'),'params_file:='+str(cfg),'autostart:=true',*args)
    def localization(self,map_path):
        cfg=self.root/'config/amcl.yaml'
        if not cfg.is_file(): raise ValueError('Missing '+str(cfg))
        self.start('map_server','ros2','run','nav2_map_server','map_server','--ros-args','-p','yaml_filename:='+str(map_path),'-p','use_sim_time:=false')
        self.start('amcl','ros2','run','nav2_amcl','amcl','--ros-args','--params-file',str(cfg))
        self.start('localization','ros2','run','nav2_lifecycle_manager','lifecycle_manager','--ros-args','-r','__node:=lifecycle_manager_localization','-p','autostart:=true','-p','node_names:=[map_server, amcl]')
    def slam(self):
        cfg=self.root/'install/motor_bridge/share/motor_bridge/config/slam.yaml'
        if not cfg.is_file(): raise ValueError('Missing '+str(cfg))
        self.start('slam','ros2','launch','slam_toolbox','online_async_launch.py','slam_params_file:='+str(cfg))
