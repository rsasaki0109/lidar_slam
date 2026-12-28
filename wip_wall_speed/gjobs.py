import yaml,json,sys
C=yaml.safe_load(open('/home/user/lidar_slam/configs/geode/rko_lio_alpha_v18.yaml'));C.update(base_frame='base_link',imu_topic='/i',lidar_topic='/l',publish_deskewed_scan=False)
C={k:v for k,v in C.items() if not k.startswith('photometric')}
s=sys.argv[1]
for n,k in (('v18',{}),('ng',dict(vehicle_stall_guard=False)),('wall',dict(wall_speed_correction=True)),('wallng',dict(wall_speed_correction=True,vehicle_stall_guard=False))):
    print(f"{s}{n} P_WALL=w_{s}{n}.txt -- {json.dumps(dict(C,**k))}")
