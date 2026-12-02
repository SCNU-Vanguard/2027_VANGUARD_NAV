#!/usr/bin/env python3
"""Manual simulation referee injector; never claims navigation success."""
import argparse
import json
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from sentry_decision_interfaces.msg import MatchState


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--namespace',default='red_standard_robot1')
    parser.add_argument('--hp',type=int,default=400)
    parser.add_argument('--ammo',type=int,default=300)
    parser.add_argument('--auto-recover',action='store_true')
    args,ros_args=parser.parse_known_args()
    rclpy.init(args=ros_args);n=Node('patrol_scenario',namespace=args.namespace)
    pub=n.create_publisher(MatchState,'decision/match_state',10)
    state={'hp':args.hp,'ammo':args.ammo,'phase':'','supply_since':None}
    def status(msg):
        data=json.loads(msg.data)
        if data['phase']!=state['phase']:
            state['phase']=data['phase'];n.get_logger().info(msg.data)
        if data['phase']=='RESUPPLY':
            state['supply_since']=state['supply_since'] or time.monotonic()
        else:state['supply_since']=None
    n.create_subscription(String,'decision/status',status,10)
    def publish():
        if args.auto_recover and state['supply_since'] and time.monotonic()-state['supply_since']>2:
            state.update(hp=400,ammo=300)
        pub.publish(MatchState(is_play=4,own_hp=state['hp'],bullet_allowance=state['ammo'],outpost_hp=1500))
    n.create_timer(.1,publish)
    try:rclpy.spin(n)
    except KeyboardInterrupt:pass
    finally:
        pub.publish(MatchState(is_play=0));n.destroy_node();rclpy.shutdown()

if __name__=='__main__':main()
