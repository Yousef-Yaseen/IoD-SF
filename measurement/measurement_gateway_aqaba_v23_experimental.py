#!/usr/bin/env python3

# ============================================================
# Framework: IoD-SF
# Case Study: Aqaba Maritime Logistics and Autonomous UAV Operations
# Version: 1.0
# Author: Yousef A. Yaseen
# Email: y.yaseen@ju.edu.jo
#
# Component: Measurement Gateway
#
# Description:
# Relays UAV positions to ns-3 and RSSI to the leader.
# ============================================================

"""Aqaba experimental Measurement VM gateway.

Data path:
  Leader relays UAV1-UAV5 positions -> Measurement OOB(192.168.0.129:5701)
  Measurement -> ns-3 host OOB(192.168.0.128:5702)
  ns-3 RSSI -> Measurement OOB(192.168.0.129:5703)
  Measurement -> Leader UAV1(10.0.0.11:5704)

No CQ is computed here. Measurement is an operational relay/audit point; the
Leader computes CQ and suitability from probes plus returned ns-3 RSSI.
"""
import argparse, csv, json, math, os, socket, time

R=6378137.0

def geodetic_to_enu(lat,lon,lat0,lon0):
    lat0r=math.radians(lat0)
    return (R*math.radians(lon-lon0)*math.cos(lat0r), R*math.radians(lat-lat0))

def bind_udp(ip,port):
    s=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET,socket.SO_REUSEADDR,1)
    s.bind((ip,port)); s.setblocking(False); return s

def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--data-ip',default='192.168.0.129')
    ap.add_argument('--oob-ip',default='192.168.0.129')
    ap.add_argument('--ns3-oob-ip',default='192.168.0.128')
    ap.add_argument('--leader-ip',default='10.0.0.11')
    ap.add_argument('--position-port',type=int,default=5701)
    ap.add_argument('--ns3-position-port',type=int,default=5702)
    ap.add_argument('--rssi-oob-port',type=int,default=5703)
    ap.add_argument('--leader-rssi-port',type=int,default=5704)
    ap.add_argument('--origin-lat',type=float,default=29.471972)
    ap.add_argument('--origin-lon',type=float,default=34.976265)
    ap.add_argument('--log',default='measurement_gateway_v23_experimental.csv')
    a=ap.parse_args()
    pos=bind_udp(a.data_ip,a.position_port); rssi=bind_udp(a.oob_ip,a.rssi_oob_port)
    tx=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
    exists=os.path.exists(a.log)
    f=open(a.log,'a',newline='',buffering=1); w=csv.writer(f)
    if not exists: w.writerow(['measurement_rx_unix_ns','direction','uav_id','source_unix_ns','x_m','y_m','z_m','rssi_dbm','samples','source_ip'])
    print(f'Position input {a.data_ip}:{a.position_port} -> ns-3 OOB {a.ns3_oob_ip}:{a.ns3_position_port}')
    print(f'RSSI input {a.oob_ip}:{a.rssi_oob_port} -> Leader {a.leader_ip}:{a.leader_rssi_port}')
    try:
        while True:
            did=False
            while True:
                try: raw,src=pos.recvfrom(4096)
                except BlockingIOError: break
                did=True
                try:
                    d=json.loads(raw); uid=int(d['uav_id']); lat=float(d['lat']); lon=float(d['lon']); z=float(d.get('alt_m',0)); ts=int(d['unix_ns'])
                    if d.get('type')!='POSITION' or uid not in (1,2,3,4,5): continue
                    x,y=geodetic_to_enu(lat,lon,a.origin_lat,a.origin_lon)
                    measurement_ns=time.time_ns()
                    out=f'POS,{uid},{ts},{measurement_ns},{x:.6f},{y:.6f},{z:.6f}'
                    tx.sendto(out.encode(),(a.ns3_oob_ip,a.ns3_position_port))
                    w.writerow([time.time_ns(),'position_to_ns3',uid,ts,x,y,z,'','',src[0]])
                except Exception as e: print('Bad position:',e)
            while True:
                try: raw,src=rssi.recvfrom(4096)
                except BlockingIOError: break
                did=True
                try:
                    text=raw.decode().strip(); parts=text.split(',')
                    if len(parts) != 6 or parts[0] != 'RSSI': continue
                    uid=int(parts[1]); ts=int(parts[2]); sim_s=float(parts[3]); val=float(parts[4]); samples=int(parts[5])
                    if uid not in (2,3,4,5): continue
                    d={'type':'RSSI','uav_id':uid,'ns3_unix_ns':ts,'ns3_sim_time_s':sim_s,'rssi_dbm':val,'samples':samples,'measurement_forward_unix_ns':time.time_ns()}
                    tx.sendto(json.dumps(d,separators=(',',':')).encode(),(a.leader_ip,a.leader_rssi_port))
                    w.writerow([time.time_ns(),'rssi_to_leader',uid,ts,'','','',val,samples,src[0]])
                except Exception as e: print('Bad RSSI:',e)
            if not did: time.sleep(0.005)
    except KeyboardInterrupt: pass
    finally: pos.close(); rssi.close(); tx.close(); f.close()
if __name__=='__main__': main()
