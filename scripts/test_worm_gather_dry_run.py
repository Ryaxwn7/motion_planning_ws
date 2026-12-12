#!/usr/bin/env python3
"""Isolated ROS group/formation dry run. Never starts hardware or a speed bridge."""
import argparse
import collections
from datetime import datetime
import json
import math
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import time
import xmlrpc.client

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/formation_host/scripts'))


def capture(folder):
    import rospy,tf2_ros
    from nav_msgs.msg import OccupancyGrid,Odometry
    rospy.init_node('worm_dry_run_snapshot',anonymous=True,disable_signals=True)
    b=tf2_ros.Buffer();listener=tf2_ros.TransformListener(b)
    m=rospy.wait_for_message('/map',OccupancyGrid,timeout=8)
    q=m.info.origin.orientation
    if abs(q.x)+abs(q.y)+abs(q.z)>1e-6 or abs(q.w-1)>1e-6:raise ValueError('Rotated map not supported')
    (folder/'map.json').write_text(json.dumps({'frame':m.header.frame_id,'width':m.info.width,'height':m.info.height,'resolution':m.info.resolution,'origin':[m.info.origin.position.x,m.info.origin.position.y],'data':list(m.data)}))
    # Connect in parallel: per-topic short wait_for_message calls can expire
    # during TCPROS registration even when an established stream is healthy.
    latest={}
    subs=[rospy.Subscriber('/robot_%d/odom'%i,Odometry,lambda msg,i=i:latest.update({i:msg}),queue_size=1,tcp_nodelay=True) for i in range(1,7)]
    # AMCL post-dates map->odom; allow overlapping TF history to accumulate.
    rospy.sleep(3.)
    result={}
    for i in range(1,7):
        try:
            if i not in latest:raise ValueError('No odometry received during parallel capture')
            tf=b.lookup_transform('map','robot_%d/base_footprint'%i,rospy.Time(0),rospy.Duration(1.5))
            age=rospy.Time.now().to_sec()-latest[i].header.stamp.to_sec()
            tf_age=rospy.Time.now().to_sec()-tf.header.stamp.to_sec()
            result[i]={'fresh':0<=age<1 and -1.2<=tf_age<1,'odom_age':age,'tf_age':tf_age,'map_xy':[tf.transform.translation.x,tf.transform.translation.y],'bridge_enabled':rospy.get_param('/robot_%d/nav_twist_bridge/enabled'%i,False)}
        except Exception as e:result[i]={'fresh':False,'reason':str(e)}
    (folder/'live_robots.json').write_text(json.dumps(result,indent=2))
    print('Live snapshot only; available:',[i for i,v in result.items() if v.get('fresh')],flush=True)


def worker(folder):
    import numpy as np
    from scipy.ndimage import distance_transform_edt,label
    import rospy,rosgraph,tf2_ros,actionlib,yaml
    from geometry_msgs.msg import PoseWithCovarianceStamped,Twist,TransformStamped
    from nav_msgs.msg import OccupancyGrid,Odometry
    from std_msgs.msg import String,UInt8
    from formation_msgs.msg import ShapeTask,RobotFormationStatus
    from move_base_msgs.msg import MoveBaseAction,MoveBaseResult
    from formation_host.group_gather_core import partition,separated_centers
    uri=os.environ['ROS_MASTER_URI']
    assert uri.startswith('http://127.0.0.1:'), 'Private loopback ROS master required'
    rospy.init_node('worm_fixture',disable_signals=True)
    snapshot=json.loads((folder/'map.json').read_text());grid=np.array(snapshot['data']).reshape(snapshot['height'],snapshot['width']);res=snapshot['resolution'];ox,oy=snapshot['origin']
    free=(grid>=0)&(grid<65);clear=(distance_transform_edt(np.pad(free,1))[1:-1,1:-1]-math.sqrt(.5))*res
    labs,count=label(clear>.30);sizes=np.bincount(labs.ravel());sizes[0]=0;component=labs==int(sizes.argmax())
    ys,xs=np.where(component & (clear>.82))
    if len(xs)<2:raise ValueError('Map lacks large free regions for the synthetic fixture')
    points=np.column_stack([xs,ys]);aa=int(np.argmax(np.linalg.norm(points-points[0],axis=1)));bb=int(np.argmax(np.linalg.norm(points-points[aa],axis=1)));a=tuple(int(v) for v in points[aa]);b=tuple(int(v) for v in points[bb])
    if math.dist(a,b)*res<2.0:raise ValueError('Map lacks two connected region centers at least 2m apart')
    anchors=[(ox+(x+.5)*res,oy+(y+.5)*res) for x,y in [a,b]]
    offsets=[(-.40,-.23),(.40,-.23),(0.,.46)]
    positions=[(cx+dx,cy+dy) for cx,cy in anchors for dx,dy in offsets]
    starts=[(int(math.floor((x-ox)/res)),int(math.floor((y-oy)/res))) for x,y in positions]
    results={'private_master':uri,'fixture':'Six SYNTHETIC robot poses on the live map snapshot; no physical hardware nodes','public_master_used_for_control':False,'planning':{},'formation':{},'passed':False}
    # Assess captured physical poses without moving them or silently snapping
    # invalid starts into free space. This readiness result is separate from
    # the synthetic six-robot algorithm/ROS integration result.
    live=json.loads((folder/'live_robots.json').read_text())
    live_ids=[int(i) for i,v in live.items() if 'map_xy' in v and v.get('fresh',True)]
    if live_ids:
        live_starts=[(int(math.floor((live[str(i)]['map_xy'][0]-ox)/res)),int(math.floor((live[str(i)]['map_xy'][1]-oy)/res))) for i in live_ids]
        try:
            centers=separated_centers(grid,res,live_starts,[list(range(len(live_ids)))],.30,.80,2.,.10,'fastest',20.)
            results['live_pose_preview']={'robot_ids':live_ids,'passed':True,'centers':[[ox+(x+.5)*res,oy+(y+.5)*res] for _,x,y in centers]}
        except ValueError as exc:results['live_pose_preview']={'robot_ids':live_ids,'passed':False,'reason':str(exc)}
    elif snapshot.get('offline'):results['live_pose_preview']={'skipped':True,'reason':'Map-file mode intentionally uses no physical robot data'}
    else:results['live_pose_preview']={'robot_ids':[],'passed':False,'reason':'No fresh physical poses captured'}
    for mode in ['fixed_sizes','kmeans']:
        started=time.monotonic();groups=partition(positions,mode,[3,3],2)
        centers=separated_centers(grid,res,starts,groups,.30,.80,2.,.10,'fastest',30.)
        distance=math.dist(centers[0][1:],centers[1][1:])*res
        assert distance>=2.;assert sorted(i for g in groups for i in g)==list(range(6))
        results['planning'][mode]={'groups':[[i+1 for i in g] for g in groups],'centers':[[ox+(x+.5)*res,oy+(y+.5)*res] for _,x,y in centers],'center_distance_m':distance,'elapsed_s':time.monotonic()-started}
    # Publish map, pose and velocity messages matching the real worm interfaces.
    map_pub=rospy.Publisher('/map',OccupancyGrid,queue_size=1,latch=True)
    m=OccupancyGrid();m.header.frame_id='map';m.info.width=snapshot['width'];m.info.height=snapshot['height'];m.info.resolution=res;m.info.origin.position.x=ox;m.info.origin.position.y=oy;m.info.origin.orientation.w=1;m.data=snapshot['data'];map_pub.publish(m)
    odpub={i:rospy.Publisher('/robot_%d/odom'%i,Odometry,queue_size=1) for i in range(1,7)}
    posepub={i:rospy.Publisher('/robot_%d/robot_pose_ekf/odom_combined'%i,PoseWithCovarianceStamped,queue_size=1) for i in range(1,7)}
    costpub={i:rospy.Publisher('/robot_%d/move_base/local_costmap/costmap'%i,OccupancyGrid,queue_size=1) for i in range(1,7)}
    tfpub=tf2_ros.TransformBroadcaster();commands=collections.defaultdict(list);statuses={};tasks=[];states=[];goals=collections.Counter();subs=[]
    def command(msg,i):commands[i].append([time.monotonic(),msg.linear.x,msg.linear.y,msg.angular.z])
    def status(msg,i):statuses[i]={'task_id':msg.task_id,'shape_active':msg.shape_active,'phase':msg.phase}
    for i in range(1,7):
        subs.append(rospy.Subscriber('/robot_%d/nav_cmd_vel'%i,Twist,lambda m,i=i:command(m,i),queue_size=20))
        subs.append(rospy.Subscriber('/robot_%d/shape_assembly/status'%i,RobotFormationStatus,lambda m,i=i:status(m,i),queue_size=1))
    subs.append(rospy.Subscriber('/shape_assembly/task',ShapeTask,lambda m:tasks.append(m),queue_size=20))
    subs.append(rospy.Subscriber('/group_gather_coordinator/state',String,lambda m:states.append(json.loads(m.data)),queue_size=10))
    servers=[]
    for i in range(1,7):
        server=actionlib.SimpleActionServer('/robot_%d/move_base'%i,MoveBaseAction,auto_start=False)
        def goal(s=server,i=i):
            s.accept_new_goal();goals[i]+=1;s.set_succeeded(MoveBaseResult())
        server.register_goal_callback(goal);server.start();servers.append(server)
    def publish(_event):
        now=rospy.Time.now();transforms=[]
        for i,(x,y) in enumerate(positions,1):
            od=Odometry();od.header.stamp=now;od.header.frame_id='map';od.child_frame_id='robot_%d/base_footprint'%i;od.pose.pose.position.x=x;od.pose.pose.position.y=y;od.pose.pose.orientation.w=1;odpub[i].publish(od)
            p=PoseWithCovarianceStamped(header=od.header,pose=od.pose);posepub[i].publish(p)
            tr=TransformStamped();tr.header.stamp=now;tr.header.frame_id='map';tr.child_frame_id=od.child_frame_id;tr.transform.translation.x=x;tr.transform.translation.y=y;tr.transform.rotation.w=1;transforms.append(tr)
            # A small obstacle-free local window is a synthetic test input.
            cm=OccupancyGrid();cm.header.stamp=now;cm.header.frame_id='map';cm.info.resolution=.1;cm.info.width=30;cm.info.height=30;cm.info.origin.position.x=x-1.5;cm.info.origin.position.y=y-1.5;cm.info.origin.orientation.w=1;cm.data=[0]*900;costpub[i].publish(cm)
        tfpub.sendTransform(transforms)
    timer=rospy.Timer(rospy.Duration(.05),publish)
    processes=[];logs=[]
    def launch(args,name):
        stream=open(folder/(name+'.log'),'w');logs.append(stream);p=subprocess.Popen(args,stdout=stream,stderr=subprocess.STDOUT,start_new_session=True);processes.append(p);return p
    def wait_for(predicate,seconds,label):
        deadline=time.monotonic()+seconds
        while time.monotonic()<deadline:
            if predicate():return
            if any(p.poll() is not None for p in processes):raise RuntimeError('Test node exited while waiting for '+label)
            time.sleep(.1)
        raise RuntimeError('Timed out waiting for '+label)
    try:
        config={'robot_ids':list(range(1,7)),'namespace_prefix':'robot_','mode':'fixed_sizes','group_sizes':[3,3],'group_count':2,'robot_radius':.33,'region_radius':.80,'region_margin':.3,'min_center_distance':2.,'planning_speed':.10,'planning_timeout':30.,'pose_timeout':1.,'mission':'fastest','shape_type':'rectangle','shape_scale':1.}
        cfg=folder/'group_config.yaml';cfg.write_text(yaml.safe_dump(config))
        import xml.etree.ElementTree as ET
        launch_root=ET.Element('launch')
        inc=ET.SubElement(launch_root,'include',file=str(ROOT/'src/formation_host/launch/group_gather.launch'));ET.SubElement(inc,'arg',name='config',value=str(cfg))
        for i in range(1,7):
            ns='robot_'+str(i);group=ET.SubElement(launch_root,'group',ns=ns)
            ET.SubElement(group,'remap',{'from':'/'+ns+'/cmd_vel','to':'/'+ns+'/nav_cmd_vel'})
            inc=ET.SubElement(group,'include',file=str(ROOT/'src/formation_robot/launch/formation_robot.launch'))
            arguments={'robot_namespace':ns,'namespace_prefix':'robot_','agent_id':str(i),'agent_number':'6','robot_ids':'[1,2,3,4,5,6]','shape_assembly_config':str(ROOT/('config/worm_robot_'+str(i)+'/shape_assembly.yaml')),'robot_odom_topic_suffix':'/robot_pose_ekf/odom_combined','shape_source':'mat','shape_type':'rectangle','shape_scale':'1.0','publish_markers':'false'}
            for key,value in arguments.items():ET.SubElement(inc,'arg',name=key,value=value)
        launch_file=folder/'fixture.launch';ET.ElementTree(launch_root).write(str(launch_file),encoding='unicode')
        launch(['roslaunch',str(launch_file)],'ros_integration')
        startpub=rospy.Publisher('/group_gather/start',UInt8,queue_size=1)
        master=rosgraph.Master('/worm_fixture')
        def consumers_ready():
            subs=master.getSystemState()[1]
            expected={'/robot_%d/%s'%(i,node) for i in range(1,7) for node in ['shape_assembly_swarm','shape_task_bridge']}
            return expected.issubset(set(dict(subs).get('/shape_assembly/task',[]))) and startpub.get_num_connections()>0
        wait_for(consumers_ready,30,'12 real task consumers')
        for mode in ['fixed_sizes','kmeans']:
            rospy.set_param('/group_gather_coordinator/mode',mode);states.clear();tasks.clear();startpub.publish(UInt8(data=1))
            wait_for(lambda:any(s.get('status') in ['preview','failed'] for s in states),40,mode+' ROS preview')
            state=next(s for s in reversed(states) if s.get('status') in ['preview','failed']);assert state['status']=='preview',state
            assert not tasks,'Preview must not dispatch formation tasks'
            results['planning'][mode]['ros_preview']=state
        # Dispatch a fixed-size task through the actual task bridges/controllers.
        rospy.set_param('/group_gather_coordinator/mode','fixed_sizes');states.clear();startpub.publish(UInt8(data=2))
        wait_for(lambda:any(s.get('status') in ['dispatched','failed'] for s in states),40,'ROS task dispatch')
        state=next(s for s in reversed(states) if s.get('status') in ['dispatched','failed']);assert state['status']=='dispatched',state
        wait_for(lambda:len(tasks)>=2 and len(goals)==6,15,'six action goals')
        # Move only virtual fixture poses into the assigned formation regions.
        for task in tasks:
            for j,rid in enumerate(task.robot_ids):
                positions[rid-1]=(task.center.position.x+offsets[j][0],task.center.position.y+offsets[j][1])
        commands.clear();wait_for(lambda:len(statuses)==6 and all(s['shape_active'] for s in statuses.values()) and all(len(commands[i])>=10 for i in range(1,7)),20,'six active formation controllers')
        for i in range(1,7):
            v=np.array(commands[i])[:,1:];speed=np.linalg.norm(v[:,:2],axis=1)
            assert np.isfinite(v).all();assert max(speed)<=.100001;assert max(abs(v[:,2]))<=.250001
            assert any(speed>.001),'No nonzero in-region formation velocity for robot '+str(i)
            resolved=rospy.get_param('/robot_%d/shape_assembly_swarm/resolved_robot_ids'%i,[])
            results['formation'][str(i)]={'messages':len(v),'nonzero':int(sum(speed>.001)),'max_speed_m_s':float(max(speed)),'max_abs_wz_rad_s':float(max(abs(v[:,2]))),'status':statuses[i],'resolved_robot_ids':resolved,'action_goals_received':goals[i]}
        pubs,subs,_=master.getSystemState();motor_topics=[(t,ns) for t,ns in pubs+subs if t.endswith('/cmd_vel')]
        assert not motor_topics, motor_topics
        results['no_physical_cmd_vel_topics']=True;results['passed']=True
    finally:
        timer.shutdown()
        for p in reversed(processes):
            if p.poll() is None:os.killpg(p.pid,signal.SIGINT)
        for p in processes:
            try:p.wait(timeout=5)
            except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL)
        for s in logs:s.close()
        (folder/'results.json').write_text(json.dumps(results,indent=2)+'\n')
    print(json.dumps(results,indent=2),flush=True)


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,default=ROOT/'analysis/worm_gather_dry_run'/datetime.now().strftime('%Y%m%d_%H%M%S'));p.add_argument('--map',dest='map_file',type=Path,help='load a map YAML directly: fully offline, no live ROS connection');p.add_argument('--master',default='http://192.168.1.100:11311',help='live snapshot master only; control tests always use an isolated loopback master');p.add_argument('--reuse-snapshot',action='store_true');p.add_argument('--capture-live',action='store_true');p.add_argument('--worker',action='store_true');args=p.parse_args();folder=args.output.resolve();folder.mkdir(parents=True,exist_ok=True)
    if args.capture_live:return capture(folder)
    if args.worker:return worker(folder)
    if args.map_file:
        import yaml
        import numpy as np
        from PIL import Image
        path=args.map_file.resolve();cfg=yaml.safe_load(path.read_text());image=Path(cfg['image'])
        if not image.is_absolute():image=path.parent/image
        origin=cfg['origin']
        if abs(float(origin[2]))>1e-6:raise ValueError('Rotated map origin is not supported')
        if cfg.get('mode','trinary')!='trinary':raise ValueError('Only trinary map YAML supported')
        pixels=np.flipud(np.array(Image.open(str(image)).convert('L'))).astype(float)
        occ=pixels/255. if cfg.get('negate',0) else (255.-pixels)/255.
        grid=np.where(occ>float(cfg['occupied_thresh']),100,np.where(occ<float(cfg['free_thresh']),0,-1))
        snap={'frame':'map','width':int(grid.shape[1]),'height':int(grid.shape[0]),'resolution':float(cfg['resolution']),'origin':[float(origin[0]),float(origin[1])],'data':grid.ravel().tolist(),'source_yaml':str(path),'offline':True}
        (folder/'map.json').write_text(json.dumps(snap));(folder/'live_robots.json').write_text('{}')
        print('Fully offline map:',path,flush=True)
    elif not args.reuse_snapshot:
        from urllib.parse import urlparse
        hostname=urlparse(args.master).hostname
        if not hostname:raise ValueError('Invalid live ROS master URI')
        class BoundedTransport(xmlrpc.client.Transport):
            def make_connection(self, host):
                conn=super().make_connection(host);conn.timeout=3.;return conn
        xmlrpc.client.ServerProxy(args.master,transport=BoundedTransport()).getPid('/worm_dryrun_probe')
        with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as route:
            route.connect((hostname,11311));local_ip=route.getsockname()[0]
        capture_env=dict(os.environ,ROS_MASTER_URI=args.master,ROS_IP=local_ip);capture_env.pop('ROS_HOSTNAME',None)
        subprocess.run([sys.executable,__file__,'--capture-live','--output',str(folder)],env=capture_env,check=True,timeout=25)
    with socket.socket() as s:s.bind(('127.0.0.1',0));port=s.getsockname()[1]
    env=dict(os.environ,ROS_MASTER_URI='http://127.0.0.1:%d'%port,ROS_IP='127.0.0.1',ROS_HOME=str(folder/'ros_home'));env.pop('ROS_HOSTNAME',None)
    log=open(folder/'private_master.log','w');master=subprocess.Popen(['rosmaster','--core','-p',str(port)],env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    try:
        for _ in range(100):
            try:
                if xmlrpc.client.ServerProxy(env['ROS_MASTER_URI']).getPid('/dryrun')[0]==1:break
            except OSError:pass
            time.sleep(.1)
        else:raise RuntimeError('Private master failed to start')
        subprocess.run([sys.executable,__file__,'--worker','--output',str(folder)],env=env,check=True)
    finally:
        if master.poll() is None:os.killpg(master.pid,signal.SIGINT)
        try:master.wait(timeout=5)
        except subprocess.TimeoutExpired:os.killpg(master.pid,signal.SIGKILL)
        log.close()

if __name__=='__main__':main()
