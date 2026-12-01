"""Stand-in for tf2_ros: static transforms shared between the calibration and evaluation scripts
through a JSON file (the original ran them as two ROS nodes)."""
import json, os
STORE = os.environ.get('TF_STORE', '/tmp/tf_static.json')

class StaticTransformBroadcaster:
    def sendTransform(self, transforms):
        out = []
        for t in transforms:
            tr, r = t.transform.translation, t.transform.rotation
            out.append({'parent': t.header.frame_id.strip('/'), 'child': t.child_frame_id.strip('/'),
                        't': [tr.x, tr.y, tr.z], 'q': [r.x, r.y, r.z, r.w]})
        json.dump(out, open(STORE, 'w'))

class Buffer:
    def __init__(self, *a): self.tf = json.load(open(STORE))
    def lookup_transform(self, target, source, time, timeout=None):
        for t in self.tf:
            if t['parent'] == source and t['child'] == target:
                return ('inverse', t)
            if t['parent'] == target and t['child'] == source:
                return ('forward', t)
        raise LookupError(f'{target} <- {source}')

class TransformListener:
    def __init__(self, buf): pass
