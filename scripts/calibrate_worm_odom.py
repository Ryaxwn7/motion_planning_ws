#!/usr/bin/env python3
"""Manual angular odometry calibration. Never publishes motion commands."""
import argparse
import csv
import json
import math
import os
import threading
import time
from datetime import datetime
from pathlib import Path

import rosgraph
import rospy
from nav_msgs.msg import Odometry

ROOT = Path(__file__).resolve().parents[1]


def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))


def correction(old, actual_deg, measured_deg):
    if not all(math.isfinite(v) for v in [old,actual_deg,measured_deg]) or old <= 0:
        raise ValueError('系数或测量值无效')
    if abs(measured_deg)<30 or abs(actual_deg)<30:
        raise ValueError('测量角度太小，请至少旋转 30°，建议 360°')
    if actual_deg*measured_deg<=0:
        raise ValueError('实际方向与里程计方向不符，请先核对符号/接线，不能用负系数掩盖')
    return old*actual_deg/measured_deg


class Recorder:
    def __init__(self, topic):
        self.lock=threading.Lock(); self.latest=None;self.rows=None
        self.sub=rospy.Subscriber(topic,Odometry,self.receive,queue_size=500,tcp_nodelay=True)

    def receive(self,msg):
        q=msg.pose.pose.orientation
        row=(time.monotonic(),msg.header.stamp.to_sec(),yaw(q),msg.twist.twist.angular.z,
             msg.pose.pose.position.x,msg.pose.pose.position.y)
        if not all(math.isfinite(x) for x in row):return
        with self.lock:
            self.latest=row
            if self.rows is not None:self.rows.append(row)

    def start(self):
        with self.lock:
            if self.latest is None or time.monotonic()-self.latest[0]>.5:
                raise ValueError('没有新鲜里程计，请先启动车端硬件并检查话题')
            if abs(self.latest[3])>.02:raise ValueError('车辆仍在旋转，请先停稳再开始')
            self.rows=[self.latest]

    def finish(self):
        with self.lock:
            rows=self.rows;self.rows=None;latest=self.latest
        if latest is None or time.monotonic()-latest[0]>.5:raise ValueError('结束时里程计已断流，本轮不计算系数')
        if abs(latest[3])>.02:raise ValueError('结束时车辆仍在旋转，本轮不计算系数；请停车后重测')
        return rows


def analyze(rows):
    if not rows or len(rows)<10:raise ValueError('有效样本不足')
    angle=0.;integral=0.;max_gap=0.;reverse=0.;last=rows[0]
    for row in rows[1:]:
        dt=row[1]-last[1]
        if dt<=0:raise ValueError('消息时间戳重复或倒退，本轮无效')
        max_gap=max(max_gap,dt,row[0]-last[0])
        delta=math.atan2(math.sin(row[2]-last[2]),math.cos(row[2]-last[2]))
        if abs(delta)>math.pi/2:raise ValueError('相邻样本姿态跳变超过 90°，本轮无效')
        angle+=delta;reverse+=abs(delta)
        integral+=.5*(row[3]+last[3])*dt
        last=row
    result={'sample_count':len(rows),'duration_s':rows[-1][1]-rows[0][1],
            'odom_angle_deg':math.degrees(angle),'twist_integral_deg':math.degrees(integral),
            'absolute_turn_deg':math.degrees(reverse),'max_gap_s':max_gap,
            'translation_m':math.hypot(rows[-1][4]-rows[0][4],rows[-1][5]-rows[0][5])}
    return result


def measure(recorder,rid,outdir):
    direction=input('方向：1 逆时针（正），2 顺时针（负），q 返回：').strip()
    if direction not in ('1','2'):return
    sign=1 if direction=='1' else -1
    key='odom_z_scale_positive' if sign>0 else 'odom_z_scale_negative'
    topic='/robot_%d/odom'%rid
    pubs=rosgraph.Master(rospy.get_name()).getSystemState()[0]
    sources=dict(pubs).get(topic,[])
    if not sources:
        raise ValueError('尚未启动底盘，%s 没有发布者。请在主菜单选 14 启动硬件，再选 3 遥控。'%topic)
    candidates=[node.rstrip('/')+'/'+key for node in sources if rospy.has_param(node.rstrip('/')+'/'+key)]
    if len(candidates)!=1:
        raise ValueError('无法唯一识别里程计驱动系数；发布者：%s，请检查驱动配置。'%sources)
    param=candidates[0]
    if rospy.get_param('/robot_%d/nav_twist_bridge/enabled'%rid,False):
        raise ValueError('自主速度输出仍开启；请先在菜单选择 3 进入键盘遥控模式，停止导航任务')
    old=float(rospy.get_param(param))
    print('\n当前 %s = %.6f'%(key,old))
    print('在地面标记起始朝向。请关闭自主速度输出，使用键盘遥控低速原地旋转。')
    input('车辆停稳后按回车开始记录；开始后去遥控窗口旋转，完成并停稳，再回到这里按回车结束：')
    recorder.start()
    print('记录中… 完成旋转、停车后按回车。')
    try:input()
    except BaseException:
        with recorder.lock:recorder.rows=None
        raise
    rows=recorder.finish(); result=analyze(rows)
    stamp=datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    folder=outdir/('worm%d'%rid);folder.mkdir(parents=True,exist_ok=True)
    csv_path=folder/(stamp+'.csv');json_path=folder/(stamp+'.json')
    with csv_path.open('w',newline='') as stream:
        writer=csv.writer(stream);writer.writerow(['receive_monotonic_s','stamp_s','yaw_rad','wz_rad_s','x_m','y_m']);writer.writerows(rows)
    result.update(robot_id=rid,parameter=key,old_scale=old,csv=str(csv_path))
    print('里程计累计转角：%.3f°；角速度积分：%.3f°；最大间隔：%.3fs'%(
          result['odom_angle_deg'],result['twist_integral_deg'],result['max_gap_s']))
    print('记录时长 %.1fs；起终点位移 %.3fm'%(result['duration_s'],result['translation_m']))
    try:
        if result['max_gap_s']>.5:raise ValueError('数据间隔超过 0.5 秒，请改善链路后重测')
        if float(rospy.get_param(param))!=old:raise ValueError('测量期间驱动系数改变，本轮无效')
        if sign*result['odom_angle_deg']<=0:raise ValueError('里程计旋转方向与选择不符')
        text=input('输入独立测量的实际旋转角度（度，填正数；完整一圈填 360）：').strip()
        actual=sign*float(text)
        if sign*actual<=0:raise ValueError('请输入正数角度')
        if result['absolute_turn_deg']>abs(result['odom_angle_deg'])*1.15+5:
            raise ValueError('存在明显反向旋转，请分开单方向测量')
        if abs(result['twist_integral_deg']-result['odom_angle_deg'])>max(5,.05*abs(result['odom_angle_deg'])):
            raise ValueError('姿态积分与角速度积分不一致，请检查时间戳和数据后重测')
        suggested=correction(old,actual,result['odom_angle_deg'])
        result.update(actual_angle_deg=actual,suggested_scale=suggested,valid=True)
        print('\n建议配置：\n%s: %.6f'%(key,suggested))
        print('只生成建议，未修改参数。修改 base_serial.launch 后重启底盘驱动才生效。')
    except (ValueError,KeyError) as exc:
        result.update(valid=False,reason=str(exc));print('本轮不输出系数：',exc)
    finally:
        json_path.write_text(json.dumps(result,indent=2,ensure_ascii=False)+'\n')
        print('测量结果：',json_path)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--robot-id',type=int,choices=[1,2,3,4,5,6])
    parser.add_argument('--output',type=Path,default=ROOT/'calibration_results')
    args=parser.parse_args()
    rid=args.robot_id or int(input('机器人编号（1～6）：'))
    if rid not in range(1,7):raise ValueError('机器人编号必须为 1～6')
    if not rosgraph.is_master_online():raise ValueError('ROS master 未连接，请先从基本测试菜单启动硬件')
    rospy.init_node('worm_odom_calibration',anonymous=True,disable_signals=True)
    recorder=Recorder('/robot_%d/odom'%rid)
    print('本程序读取原始轮式 /robot_%d/odom；实际角度请用地面标记等独立测量，不使用 AMCL/EKF 当真值。'%rid)
    while not rospy.is_shutdown():
        try:measure(recorder,rid,args.output)
        except ValueError as exc:print('无法测量：',exc)
        if input('回车继续下一轮，q 退出：').strip().lower()=='q':break

if __name__=='__main__':
    try:main()
    except KeyboardInterrupt:print('\n已退出；本程序不控制底盘，请在遥控窗口确认停车。')
    except (ValueError,rospy.ROSException) as exc:raise SystemExit(str(exc))
