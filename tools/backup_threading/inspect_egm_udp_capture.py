"""Offline analyzer for Wireshark loopback EGM capture (*.pcapng).

Requires Wireshark/TShark installed on Windows and the project's src/egm_pb2.py.
Only READS a recorded file. Does not send packets or control the robot.

UDP capture timestamps are OS capture timestamps, NOT proof ABB consumed a
specific correction at that instant. 'planned' is processed controller output.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import shutil
import statistics
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))


def tshark_binary():
    candidate = shutil.which('tshark')
    if candidate:
        return candidate
    if sys.platform == 'win32':
        location = Path(r'C:\Program Files\Wireshark\tshark.exe')
        if location.is_file():
            return str(location)
    raise SystemExit('TShark not found. Install Wireshark with Npcap and TShark, or add tshark.exe to PATH.')


def sfield(obj, name):
    try:
        return getattr(obj, name) if obj.HasField(name) else None
    except (ValueError, AttributeError):
        return None


def pxyz(obj):
    cart = sfield(obj,'cartesian')
    p = sfield(cart,'pos') if cart is not None else None
    return (p.x,p.y,p.z) if p is not None else (None,None,None)


def summarize(values):
    if not values:
        return {'n':0,'median':None,'p95':None,'max':None}
    values.sort()
    return {'n':len(values), 'median':statistics.median(values),
            'p95':values[min(len(values)-1,math.ceil(len(values)*.95)-1)],
            'max':values[-1]}


def main():
    parser=argparse.ArgumentParser(description='Decode EGM UDP packets from pcapng; NO robot commands.')
    parser.add_argument('pcap',help='Wireshark .pcapng from localhost adapter with UDP port 6510')
    parser.add_argument('--out',default='',help='Output packet CSV; default next to pcap')
    args=parser.parse_args()
    src=Path(args.pcap)
    if not src.is_file():
        parser.error(f'Capture not found: {src}')
    dest=Path(args.out or str(src.with_name(src.stem+'_EGM_decoded.csv')))
    dest.parent.mkdir(parents=True,exist_ok=True)
    try:
        from src import egm_pb2
    except Exception as exc:
        raise SystemExit(f'Cannot import src.egm_pb2: {exc}; run from project root.')
    fields=['frame.time_epoch','udp.srcport','udp.dstport','udp.payload']
    cmd=[tshark_binary(),'-n','-r',str(src),'-Y','udp.port == 6510',
         '-T','fields','-E','separator=/t','-E','quote=n']
    for f in fields:
        cmd.extend(['-e',f])
    print('Reading TShark capture (offline):',src)
    result=subprocess.run(cmd,stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True,encoding='utf-8',errors='replace')
    if result.returncode:
        raise SystemExit('TShark failed: '+result.stderr[-1500:])
    cols=['capture_epoch_s','direction','src_port','dst_port','seqno',
          'ref_x_mm','ref_y_mm','ref_z_mm','abb_planned_x_mm','abb_planned_y_mm','abb_planned_z_mm',
          'capture_interval_ms','ref_delta_mm','abb_header_tm_ms']
    packet_counts={'python_to_abb':0,'abb_to_python':0}
    payload_missing=0; parse_errors=0
    last_time={};last_pos={};last_seq={};seq_discontinuities={};gaps={key:[] for key in packet_counts}
    records=[]
    for line in result.stdout.splitlines():
        parts=line.split('\t')
        if len(parts)<4:
            continue
        try:
            t=float(parts[0]); src_port=int(parts[1]); dst_port=int(parts[2]);
        except ValueError:
            continue
        if src_port==6510:
            direction='python_to_abb'
        elif dst_port==6510:
            direction='abb_to_python'
        else:
            continue
        hexdata=parts[3].replace(':','').strip()
        if not hexdata:
            payload_missing+=1
            continue
        try:
            binary=bytes.fromhex(hexdata)
            message=egm_pb2.EgmSensor() if direction=='python_to_abb' else egm_pb2.EgmRobot()
            message.ParseFromString(binary)
            header=sfield(message,'header')
            if header is None or not header.HasField('seqno'):
                parse_errors+=1;continue
            seqno=int(header.seqno)
            if direction=='python_to_abb':
                planned=sfield(message,'planned');ref=pxyz(planned) if planned is not None else (None,)*3
                abc=(None,)*3
            else:
                ref=(None,)*3
                planned=sfield(message,'planned');abc=pxyz(planned) if planned is not None else (None,)*3
            dt=(t-last_time[direction])*1000 if direction in last_time else None
            delta=None
            if ref[0] is not None and direction in last_pos:
                delta=math.dist(ref,last_pos[direction])
            row={'capture_epoch_s':t,'direction':direction,'src_port':src_port,'dst_port':dst_port,
                 'seqno':seqno,'ref_x_mm':ref[0],'ref_y_mm':ref[1],'ref_z_mm':ref[2],
                 'abb_planned_x_mm':abc[0],'abb_planned_y_mm':abc[1],'abb_planned_z_mm':abc[2],
                 'capture_interval_ms':dt,'ref_delta_mm':delta,
                 'abb_header_tm_ms':int(header.tm) if header.HasField('tm') else None}
            records.append(row)
            packet_counts[direction]+=1
            if dt is not None:
                gaps[direction].append(dt)
            if direction in last_seq and seqno-last_seq[direction]!=1:
                seq_discontinuities[direction]=seq_discontinuities.get(direction,0)+1
            last_seq[direction]=seqno
            if ref[0] is not None:
                last_pos[direction]=ref
            last_time[direction]=t
        except Exception:
            parse_errors+=1
            continue
    with dest.open('w',newline='',encoding='utf-8') as f:
        writer=csv.DictWriter(f,fieldnames=cols);writer.writeheader();writer.writerows(records)
    summary={
        'capture':str(src),'output':str(dest),'packets_parsed':packet_counts,
        'payload_missing':payload_missing,'parse_errors':parse_errors,
        'sequence_discontinuity_counts':seq_discontinuities,
        'interval_ms':{key:summarize(gaps[key]) for key in gaps},
        'capture_time_note':'Windows/Npcap packet timestamps are NOT ABB correction-consumption timestamps.',
        'abb_planned_note':'EgmRobot.planned is controller planned output, not raw received packet acknowledgement.',
    }
    sumfile=dest.with_name(dest.stem+'_summary.json')
    sumfile.write_text(json.dumps(summary,indent=2,ensure_ascii=False)+'\n',encoding='utf-8')
    print('Decoded packets:',packet_counts)
    print('Interval ms:',summary['interval_ms'])
    print('Packet CSV:',dest)
    print('Summary:',sumfile)

if __name__=='__main__':
    main()
