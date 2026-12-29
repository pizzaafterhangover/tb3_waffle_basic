import math, sys, time, numpy as np, rclpy
from rclpy.qos import qos_profile_sensor_data as Q, QoSProfile, DurabilityPolicy
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener
rclpy.init(); n=rclpy.create_node('look_only_gap'); g={}; S=[]
T=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
for k,t in(('map','/map'),('glob','/global_costmap/costmap'),('loc','/local_costmap/costmap')): n.create_subscription(OccupancyGrid,t,lambda m,k=k:g.__setitem__(k,m),T)
n.create_subscription(LaserScan,'/scan',S.append,Q); b=Buffer(); TransformListener(b,n); t=time.time()
while time.time()-t<4: rclpy.spin_once(n,timeout_sec=.05)
o={}; yaw=lambda q: math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
for k,m in g.items(): o[k]=np.array(m.data,dtype=np.int16).reshape(m.info.height,m.info.width); o[k+'_i']=[m.info.resolution,m.info.origin.position.x,m.info.origin.position.y]
for f in('base_footprint','odom'): p=b.lookup_transform('map',f,rclpy.time.Time()).transform; o['tf_'+f]=[p.translation.x,p.translation.y,yaw(p.rotation)]
o['r']=np.array(S[-1].ranges); o['a']=[S[-1].angle_min,S[-1].angle_increment,S[-1].range_min,S[-1].range_max]
np.savez_compressed(sys.argv[1],**o); print('got',sorted(o),len(S))
