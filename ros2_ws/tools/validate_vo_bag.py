#!/usr/bin/env python3
"""Read every compressed message and check reference RGB-D/timing completeness."""
import argparse
from collections import Counter,defaultdict
import hashlib
import json
from pathlib import Path
import struct

from rclpy.serialization import deserialize_message
import rosbag2_py
from sensor_msgs.msg import CameraInfo,Image
from tf2_msgs.msg import TFMessage
import yaml

CAMERA = ['/camera/color/image_raw','/camera/aligned_depth_to_color/image_raw',
          '/camera/color/camera_info','/camera/aligned_depth_to_color/camera_info']


def header(data):
    endian = '<' if data[1]&1 else '>'
    seconds,nanos,length = struct.unpack_from(endian+'iII',data,4)
    frame = data[16:16+length-1].decode()
    return seconds*1_000_000_000+nanos,frame


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag',type=Path)
    parser.add_argument('--output',required=True,type=Path)
    args = parser.parse_args()
    info = yaml.safe_load((args.bag/'metadata.yaml').read_text())['rosbag2_bagfile_information']
    expected = {t['topic_metadata']['name']:t['message_count'] for t in info['topics_with_message_count']}
    reader = rosbag2_py.SequentialCompressionReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(args.bag),storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('cdr','cdr'))
    counts,stamps,frames = Counter(),defaultdict(set),defaultdict(set)
    static_edges = set()
    examples = {}
    maximum_camera_receipt_delay_ns = 0
    while reader.has_next():
        topic,data,receipt = reader.read_next()
        counts[topic] += 1
        if topic in CAMERA:
            stamp,frame = header(data)
            stamps[topic].add(stamp);frames[topic].add(frame)
            maximum_camera_receipt_delay_ns = max(maximum_camera_receipt_delay_ns,abs(receipt-stamp))
            if topic not in examples:
                cls = CameraInfo if topic.endswith('camera_info') else Image
                message = deserialize_message(data,cls)
                example = {'width':message.width,'height':message.height,'frame_id':message.header.frame_id}
                if cls is Image:example['encoding']=message.encoding
                else:example['k']=list(message.k)
                examples[topic]=example
        elif topic == '/tf_static':
            message = deserialize_message(data,TFMessage)
            static_edges.update((t.header.frame_id,t.child_frame_id) for t in message.transforms)
    del reader
    assert dict(counts)==expected,'Metadata/message counts differ'
    required = [*CAMERA,'/tf_static','/tf','/clock','/vo/odom','/vo/odom_info',
                '/ground_truth/odometry','/cmd_vel']
    assert all(counts[topic]>0 for topic in required),'Missing required recorded topics'
    assert all(frames[topic]=={'camera_color_optical_frame'} for topic in CAMERA)
    begin = max(min(stamps[topic]) for topic in CAMERA)
    end = min(max(stamps[topic]) for topic in CAMERA)
    interior = [{stamp for stamp in stamps[topic] if begin<=stamp<=end} for topic in CAMERA]
    assert all(values==interior[0] for values in interior),'RGB-D/CameraInfo messages missing in common interval'
    assert len(interior[0])>=8
    assert maximum_camera_receipt_delay_ns<1_000_000_000,'Bag timestamps are not simulated sensor times'
    assert ('base_footprint','base_link') in static_edges
    assert any(child=='camera_color_optical_frame' for _,child in static_edges)
    assert all('world' not in edge and 'map' not in edge for edge in static_edges)
    assert {v['width'] for v in examples.values()}=={640} and {v['height'] for v in examples.values()}=={480}
    assert examples[CAMERA[0]]['encoding']=='rgb8' and examples[CAMERA[1]]['encoding']=='32FC1'
    assert examples[CAMERA[2]]['k']==examples[CAMERA[3]]['k']
    paths = [args.bag/path for path in info['relative_file_paths']]
    def digest(path):
        value = hashlib.sha256()
        with path.open('rb') as stream:
            for chunk in iter(lambda:stream.read(4*1024*1024),b''):value.update(chunk)
        return value.hexdigest()
    report = {'status':'PASS','bag':str(args.bag),'all_messages_read_and_decompressed':True,
              'message_counts':dict(counts),'synchronized_rgbd_frames':len(interior[0]),
              'camera_max_abs_receipt_header_delta_ms':maximum_camera_receipt_delay_ns/1e6,
              'compression_mode':info['compression_mode'],'compression_format':info['compression_format'],
              'camera_examples':examples,'static_tf_edges':sorted([list(edge) for edge in static_edges]),
              'storage_bytes':sum(p.stat().st_size for p in paths),
              'sha256':{p.name:digest(p) for p in paths}}
    args.output.write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2),flush=True)


if __name__ == '__main__':
    main()
